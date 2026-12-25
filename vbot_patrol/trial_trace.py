"""Review a timestamped field trace. No robot communication or route export."""

import argparse
import json
import math
import re

from field import ROOT, save


def point(p):
    return p["x"], p["y"]


def gap(a, b):
    return math.dist(point(a), point(b))


def heading(a, b):
    return math.degrees(math.atan2(b["y"] - a["y"], b["x"] - a["x"]))


def error(p, a, b):
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    x, y = p["x"] - a["x"], p["y"] - a["y"]
    n = dx * dx + dy * dy
    t = max(0, min(1, (x * dx + y * dy) / n)) if n else 0
    return math.hypot(x - t * dx, y - t * dy)


def deviation(pts, i, j):
    return max((error(p, pts[i], pts[j]) for p in pts[i + 1 : j]), default=0.0)


def turn(a, p, b):
    return math.remainder(heading(p, b) - heading(a, p), 360)


def sparse(pts, tolerance, limit=6.0):
    """Shortest subsequence within chord tolerance. No interpolation across turns."""
    n = len(pts)
    best = {0: (0, 0.0, -1)}
    for j in range(1, n):
        if j < n - 1 and pts[j]["observed_speed_m_s"] < 0.12:
            continue
        for i, (num, cost, _) in list(best.items()):
            d = gap(pts[i], pts[j])
            if not 0.35 <= d <= limit:
                continue
            e = deviation(pts, i, j)
            if e > tolerance:
                continue
            score = (num + 1, cost + e * e, i)
            if j not in best or score < best[j]:
                best[j] = score
    if n - 1 not in best:
        raise ValueError("无法在给定弦误差和间距内提取轨迹，请人工核查")
    ids = [n - 1]
    while ids[-1]:
        ids.append(best[ids[-1]][2])
    return ids[::-1]


def sample(row):
    s = row["s"]
    return dict(
        x=s["x"],
        y=s["y"],
        yaw=math.degrees(s["yaw"]),
        stamp=s["stamp"],
        distance=row["distance"],
        keyframes=s["keyframes"],
        observed_speed_m_s=s["speed"],
        origin="trajectory",
        verified=False,
    )


def eligible(row):
    s = row["s"]
    return (
        row["tracking"]
        and row["posture"] == "站立"
        and row["system_ok"]
        and row["imu"]
        and not row["interrupted"]
        and s["lidar"] >= 100
        and not s["fault"]
        and not s["charging"]
    )


def review(doc, rows):
    binding = doc["binding"]
    marks = [dict(p, origin="survey", verified=False) for p in doc["points"]]
    ids = [p["id"] for p in marks]
    if (
        doc["source"] != "mapping-draft"
        or len(set(ids)) != len(ids)
        or not ids
        or ids[0] != "S"
        or ids[-1] != "END"
    ):
        raise ValueError("需要同一轮完整的建图采点草稿")
    if not rows or any(
        (
            r["segment"],
            r["s"]["seq"],
            r["s"]["mode"],
            r["s"]["map_status"],
            r["s"]["odom"],
            r["s"]["map"],
            r["ip"],
        )
        != (binding["segment"], binding["seq"], 2, 1, 2, "", doc["ip"])
        for r in rows
    ):
        raise ValueError("数据中混入其他会话或地图")
    measurements = [sample(r) for r in rows if eligible(r)]
    if any(
        not all(math.isfinite(p[k]) for k in ("x", "y", "yaw", "stamp", "distance"))
        for p in measurements + marks
    ):
        raise ValueError("位置样本无效")
    if any(
        b["stamp"] <= a["stamp"] or b["distance"] < a["distance"]
        for seq in (marks, measurements)
        for a, b in zip(seq, seq[1:])
    ):
        raise ValueError("时序或里程异常")
    observed = {p["stamp"]: p for p in measurements}
    for m in marks:
        if m["stamp"] not in observed or gap(m, observed[m["stamp"]]) > 0.15:
            raise ValueError("采点时间或位置无法复核 " + m["id"])
    steps = [marks[0]]
    segments = []
    r2 = None
    serial = 0
    for start, end in zip(marks, marks[1:]):
        a, b = start["id"], end["id"]
        raw = (
            [start]
            + [p for p in measurements if start["stamp"] < p["stamp"] < end["stamp"]]
            + [end]
        )
        if len(raw) < 3:
            raise ValueError("原始样本不足")
        eps = 0.10 if a == "ROAD" else (0.20 if a == "PASS" else 0.16)
        # Pin the exit for inspection even if the side passage is nearly straight.
        cuts = [0, len(raw) - 1]
        if a == "PASS" and end["distance"] - start["distance"] > 3:
            moving = [
                i for i in range(1, len(raw) - 1) if raw[i]["observed_speed_m_s"] > 0.12
            ]
            if moving:
                cuts.insert(
                    1,
                    min(
                        moving,
                        key=lambda i: abs(raw[i]["distance"] - start["distance"] - 1.5),
                    ),
                )
        keep = [0]
        for i, j in zip(cuts, cuts[1:]):
            keep.extend(i + k for k in sparse(raw[i : j + 1], eps)[1:])
        selected = [start]
        for idx in keep[1:-1]:
            serial += 1
            label = "绕障出口候选" if idx in cuts else "轨迹途经候选"
            selected.append(dict(raw[idx], id=f"V-T{serial:03d}", label=label))
        selected.append(end)
        bends = []
        for p, q, r in zip(selected, selected[1:], selected[2:]):
            change = round(turn(p, q, r), 2)
            bends.append(dict(id=q["id"], turn_deg=change))
        if (a, b) == ("P3", "BIN2") and "R2" not in ids and bends:
            angle = min(bends, key=lambda t: t["turn_deg"])
            if angle["turn_deg"] < -15:
                candidate = next(p for p in selected if p["id"] == angle["id"])
                candidate["label"] = "右转弯 R2 候选，未独立采点"
                r2 = dict(candidate, turn_deg=angle["turn_deg"])
        steps.extend(selected[1:])
        gaps = [
            dict(
                start_stamp=p["stamp"],
                end_stamp=q["stamp"],
                duration_s=round(q["stamp"] - p["stamp"], 3),
                displacement_m=round(gap(p, q), 3),
                distance=q["distance"],
            )
            for p, q in zip(raw, raw[1:])
            if q["stamp"] - p["stamp"] > 1.45 or gap(p, q) > 0.6
        ]
        segments.append(
            {
                "from": a,
                "to": b,
                "recorded_m": round(end["distance"] - start["distance"], 3),
                "displacement_m": round(gap(start, end), 3),
                "bearing_deg": round(heading(start, end), 2),
                "heading_change_deg": round(
                    math.remainder(end["yaw"] - start["yaw"], 360), 2
                ),
                "unrefined_error_m": round(deviation(raw, 0, len(raw) - 1), 4),
                "tolerance_m": eps,
                "max_error_m": round(
                    max(deviation(raw, i, j) for i, j in zip(keep, keep[1:])), 4
                ),
                "max_step_m": round(
                    max(gap(p, q) for p, q in zip(selected, selected[1:])), 3
                ),
                "bends": bends,
                "gaps": gaps,
                "samples": len(raw),
            }
        )
    return dict(
        source="trial-trace-review",
        map=doc["map"],
        binding=binding,
        verified=False,
        missing=[key for key in ("R2", "P5") if key not in ids],
        r2_candidate=r2,
        note="仅离线核对，不能用于发车。机头朝向和折线转角为度，右转为负。弦误差仅针对有效样本。缺测段、转弯和绕障净空须实地核验。",
        steps=steps,
        segments=segments,
    )


def build(name, root=ROOT):
    if not re.fullmatch("[A-Za-z0-9_-]{1,64}", name):
        raise ValueError("地图名无效")
    doc = json.loads(
        (root / "surveys" / (name + "_mapping") / "points.partial").read_text()
    )
    if doc["map"] != name:
        raise ValueError("地图名不符")
    with (root / "maps" / name / "mapping_poses.jsonl").open() as f:
        data = review(doc, [json.loads(line) for line in f])
    path = root / "surveys" / (name + "_return") / "path_review.json"
    save(path, data)
    return path, data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", required=True)
    path, data = build(parser.parse_args().map)
    print(path, "离线草稿", len(data["steps"]), "个点，未独立采集", data["missing"])
    print("R2 候选", data["r2_candidate"])
    for s in data["segments"]:
        print(
            s["from"],
            s["to"],
            "位移",
            s["displacement_m"],
            "米 机头变化",
            s["heading_change_deg"],
            "度 弦误差",
            s["unrefined_error_m"],
            "→",
            s["max_error_m"],
            "米 缺口",
            len(s["gaps"]),
        )
