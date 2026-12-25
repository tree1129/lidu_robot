"""Extract unlabelled stops from a single recorded mapping run, offline only."""

import argparse
import json
import math
import re
from collections import deque
from datetime import datetime

from field import ROOT, save
from site_survey import measure


def stationary(row, run):
    s = row["s"]
    return (
        row["segment"] == run["segment"]
        and s["seq"] == run["seq"]
        and s["stamp"] >= run["stamp"]
        and (s["mode"], s["map_status"], s["odom"]) == (2, 1, 2)
        and not s["map"]
        and s["loc"] not in (4, 6)
        and row["tracking"]
        and not row["interrupted"]
        and row["system_ok"]
        and row["imu"]
        and row["posture"] == "站立"
        and not s["charging"]
        and not s["fault"]
        and s["lidar"] >= 100
        and 0 <= s["speed"] <= 0.08
        and abs(s["turn"]) <= 0.12
        and all(math.isfinite(s[k]) for k in ("x", "y", "yaw", "stamp"))
        and math.isfinite(row["distance"])
    )


def local(stamp):
    return datetime.fromtimestamp(stamp).astimezone().isoformat(timespec="milliseconds")


def pauses(lines, run):
    recent = deque(maxlen=6)
    stops = []
    active = None
    for line_no, line in enumerate(lines, 1):
        try:
            row = json.loads(line)
            if not stationary(row, run):
                recent.clear()
                active = None
                continue
            s = row["s"]
            recent.append(dict(s, line=line_no, distance=row["distance"]))
        except (KeyError, TypeError, ValueError):
            # Input can be concurrently appended. Never join across a bad record.
            recent.clear()
            active = None
            continue
        try:
            pose = measure(recent)
        except ValueError:
            active = None
            continue
        if active and (
            math.hypot(pose["x"] - active["x"], pose["y"] - active["y"]) > 0.15
            or abs(math.remainder(pose["yaw"] - active["yaw"], 360)) > 8
        ):
            # A slow creep can pass each short window. Start an independent sample.
            recent.clear()
            active = None
            continue
        if not active:
            first = recent[0]
            active = dict(
                start_local=local(first["stamp"]),
                start_stamp=first["stamp"],
                start_distance=first["distance"],
                first_line=first["line"],
                samples=list(recent),
                **pose,
            )
            stops.append(active)
        active.update(
            end_local=local(s["stamp"]),
            end_stamp=s["stamp"],
            end_distance=row["distance"],
            last_line=line_no,
            count=line_no - active["first_line"] + 1,
        )
    return stops


def extract(name, root=ROOT):
    if not re.fullmatch("[A-Za-z0-9_-]{1,64}", name):
        raise ValueError("地图名不合法")
    run = json.loads((root / "maps" / name / "mapping_session.json").read_text())
    if run["suggested_map_name"] != name:
        raise ValueError("地图会话不匹配")
    log = (root / run["session"] / "poses.jsonl").resolve()
    if log.parent.parent != (root / "survey-log").resolve():
        raise ValueError("轨迹文件路径无效")
    with log.open("rb") as stream:
        stops = pauses(stream, run)
    out = root / "surveys" / (name + "_mapping") / "pauses.json"
    save(
        out,
        dict(
            source="mapping-pause-candidates",
            map=name,
            log=str(log.relative_to(root.resolve())),
            segment=run["segment"],
            seq=run["seq"],
            stamp=run["stamp"],
            note="仅供人工补标。位置为首个连续六帧的中值，朝向为圆均值（度），原始样本朝向为弧度。时间取机载时间戳并转换为本地时间。未校验，不用于导航。",
            pauses=stops,
        ),
    )
    return out, stops


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="从本机轨迹提取建图期间的停稳候选")
    parser.add_argument("--map", required=True)
    path, stops = extract(parser.parse_args().map)
    print(f"共 {len(stops)} 处候选，待人工核对。{path}")
    for p in stops:
        print(
            f"{p['start_local']} ～ {p['end_local']}  里程 {p['start_distance']:.2f} m"
            f"  X {p['x']:.3f}  Y {p['y']:.3f}  朝向 {p['yaw']:.2f}°  {p['count']} 帧"
        )
