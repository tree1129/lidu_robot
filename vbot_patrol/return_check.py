#!/usr/bin/env python3
"""Offline return-leg checks. No robot connection and no motion authorization."""

import argparse
import json
import math
import os
import re
import tempfile
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
TZ = timezone(timedelta(hours=8))
GAP = 1.5
NOTE = "只读历史记录。近轨迹不能代替坐标核验。返程方向与采点朝向可不同，停留期间的样本也计入全样本统计。"


def read(p):
    return json.loads(p.read_text(encoding="utf8"))


def stream(p):
    with p.open("rb") as f:
        for line in f:
            if line.endswith(b"\n"):
                yield json.loads(line)


def wall(t):
    return datetime.fromtimestamp(t, TZ).isoformat(timespec="milliseconds")


def pt(s):
    return s["x"], s["y"]


def distribution(numbers):
    values = sorted(numbers)
    if not values:
        return None
    return {
        key: round(values[math.ceil(len(values) * q) - 1], 3)
        for key, q in (("p50", 0.5), ("p90", 0.9), ("p95", 0.95), ("max", 1))
    }


def segments(rows, run):
    prev = None
    for r in rows:
        s = r["s"]
        if not (
            r["segment"] == run["segment"]
            and s["seq"] == run["seq"]
            and s["mode"] == 2
            and s["odom"] == 2
            and r["tracking"]
        ):
            prev = None
            continue
        if prev and 0 < s["stamp"] - prev["stamp"] <= GAP:
            dx, dy = s["x"] - prev["x"], s["y"] - prev["y"]
            l2 = dx * dx + dy * dy
            if 0 < l2 <= 1:
                yield prev["x"], prev["y"], dx, dy, l2
        prev = s


def nearest(s, lines):
    x, y = pt(s)
    best = math.inf
    for a, b, u, v, l2 in lines:
        dx, dy = x - a, y - b
        if abs(dx) > 1 + best or abs(dy) > 1 + best:
            continue
        k = min(1, max(0, (dx * u + dy * v) / l2))
        best = min(best, math.hypot(dx - k * u, dy - k * v))
    return best


def offset(s, p):
    yaw = math.degrees(s["yaw"])
    return {
        "distance_m": round(math.dist(pt(s), pt(p)), 3),
        "yaw_deg": round(yaw, 2),
        "delta_deg": round(math.remainder(yaw - p["yaw"], 360), 2),
        "planned_deg": p["yaw"],
        "xy_m": list(pt(s)),
        "time": wall(s["stamp"]),
        "stamp": s["stamp"],
    }


def analyze(rows, name, seq, segment, start, lines, points, now):
    if not lines:
        raise ValueError("无有效参照轨迹")
    intervals = []
    gaps = []
    valid = []
    dists = []
    moving = []
    deltas = []
    duplicates = backwards = 0
    prior = None
    latest = None
    last_received = None
    seen = set()
    for r in rows:
        s = r["s"]
        t = s["stamp"]
        if t < start and prior is None:
            continue
        dt = t - prior["s"]["stamp"] if prior else None
        if dt is not None:
            if dt > 0:
                deltas.append(dt)
                if dt > GAP:
                    gaps.append(
                        {"start": wall(t - dt), "end": wall(t), "seconds": round(dt, 3)}
                    )
            if dt < 0:
                backwards += 1
        if t in seen:
            duplicates += 1
        if s["map"] != name or s["seq"] != seq or r["segment"] != segment:
            state = "参考系或地图改变"
        elif s["mode"] != 3 or s["loc"] != 3 or s["map_status"] != 4:
            state = "未定位"
        elif (
            s["odom"] != 2
            or not r["tracking"]
            or r["interrupted"]
            or not r["imu"]
            or s["lidar"] < 100
        ):
            state = "传感跟踪异常"
        elif (
            t in seen
            or (dt is not None and dt <= 0)
            or (
                prior
                and (
                    r["odom_stamp"] <= prior["odom_stamp"]
                    or r["lidar_stamp"] <= prior["lidar_stamp"]
                )
            )
        ):
            state = "时间戳未推进"
        elif not all(math.isfinite(s[k]) for k in ("x", "y", "yaw", "speed")):
            state = "位姿异常"
        else:
            state = "有效"
        seen.add(t)
        if (
            not intervals
            or intervals[-1]["state"] != state
            or (dt is not None and dt > GAP)
        ):
            intervals.append({"state": state, "start": wall(t), "samples": 0})
        intervals[-1].update(end=wall(t), samples=intervals[-1]["samples"] + 1)
        latest = state
        prior = r
        last_received = r["received"]
        if state == "有效":
            valid.append(s)
            d = nearest(s, lines)
            dists.append(d)
            if s["speed"] > 0.08:
                moving.append(d)
    if not prior:
        raise ValueError("尚无本轮返程记录")
    nearest_pts = (
        {
            p["id"]: offset(min(valid, key=lambda s: math.dist(pt(s), pt(p))), p)
            for p in points
        }
        if valid
        else {}
    )
    origin = next(p for p in points if p["id"] == "S")
    current = offset(prior["s"], origin) if latest == "有效" else None
    if now is None:
        now = time.time()
    age = round(now - last_received, 2)
    return {
        "map": name,
        "generated_at": wall(now),
        "start": wall(start),
        "latest": latest,
        "age_s": age,
        "stale": not 0 <= age < 2.6,
        "last_sample": wall(prior["s"]["stamp"]),
        "standing": prior.get("posture") == "站立",
        "stable": prior.get("stable", False),
        "samples": sum(i["samples"] for i in intervals),
        "valid": len(valid),
        "moving_samples": len(moving),
        "lost_intervals": [i for i in intervals if i["state"] != "有效"],
        "intervals": intervals,
        "duplicates": duplicates,
        "backwards": backwards,
        "interval_seconds": distribution(deltas),
        "gaps": gaps,
        "gap_threshold_s": GAP,
        "distance_to_track_m": distribution(dists),
        "moving_distance_to_track_m": distribution(moving),
        "waypoint_nearest": nearest_pts,
        "current_from_start": current,
        "note": NOTE,
    }


def report(name, root=ROOT):
    if not re.fullmatch("[A-Za-z0-9_-]{1,64}", name):
        raise ValueError("地图名错误")
    folder = root / "maps" / name
    cfg = read(folder / "mapping_session.json")
    ref = read(folder / "relocalization_end.json")
    doc = read(root / "surveys" / (name + "_mapping") / "points.partial")
    if not (
        cfg["suggested_map_name"] == doc["map"] == ref["map"] == name
        and ref["tracking_confirmed"]
        and ref["odom_seq"] == cfg["seq"]
    ):
        raise ValueError("地图与参考记录不匹配")
    log = (root / cfg["session"] / "poses.jsonl").resolve()
    if log.parent.parent != (root / "survey-log").resolve():
        raise ValueError("轨迹路径无效")
    start = next(e["stamp"] for e in ref["direct_slam_events"] if e["loc_status"] == 3)
    segment = next(
        r["segment"]
        for r in ref["readings"]
        if r["s"]["stamp"] >= start and r["s"]["loc"] == 3
    )
    data = analyze(
        stream(log),
        name,
        ref["odom_seq"],
        segment,
        start,
        list(segments(stream(folder / "mapping_poses.jsonl"), cfg)),
        doc["points"],
        None,
    )
    out = root / "surveys" / (name + "_return") / "summary.json"
    out.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.NamedTemporaryFile(
        mode="w", encoding="utf8", dir=out.parent, delete=False
    ) as f:
        json.dump(data, f, ensure_ascii=False, indent=2, allow_nan=False)
    os.replace(f.name, out)
    return data, out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", required=True)
    r, out = report(parser.parse_args().map)
    print(
        f"{r['last_sample']}　{r['latest']}（{'日志过期' if r['stale'] else '采样正常'}） 有效 {r['valid']}/{r['samples']}  异常段 {len(r['lost_intervals'])}  重复 {r['duplicates']}  倒序 {r['backwards']}  间断 {len(r['gaps'])}"
    )
    print(
        "移动时最近轨迹距离（米）",
        r["moving_distance_to_track_m"],
        "采样间隔（秒）",
        r["interval_seconds"],
    )
    c = r["current_from_start"]
    if c:
        print(
            f"末帧距起点 {c['distance_m']} 米，朝向偏差 {c['delta_deg']}°，停稳 {r['stable']}"
        )
    print(
        "途经点最近距离（米）",
        " ".join(
            f"{k} {v['distance_m']:.2f}" for k, v in r["waypoint_nearest"].items()
        ),
    )
    print(NOTE, out)
