"""Merge a localized return stop with the independent outbound survey. No robot I/O."""

import json
import math
import shutil

from field import ROOT, save
from route import estimate, located
from trial_trace import error, gap, heading, review

RENUMBER = {"P3": "P4", "P4": "P5"}
ORDER5 = "S R1 P1 P2 BIN1 BIKE P3 FIRE ROAD PASS P4 BIN2 GREEN P5 END".split()


def fuse(trace, fix):
    from copy import deepcopy

    t = deepcopy(trace)
    b = t["binding"]
    rows = fix["samples"]
    p = fix["point"]
    if (
        fix["source"] != "return-localized"
        or fix["map"] != t["map"]
        or fix["binding"] != dict(log=b["log"], seq=b["seq"], segment=b["segment"] + 1)
        or p["id"] != "P3"
        or p["verified"] is not False
        or len(rows) != 10
        or t["missing"] != ["R2", "P5"]
    ):
        raise ValueError("补点采集的地图或会话不符")
    ss = [r["s"] for r in rows]
    for r, s in zip(rows, ss):
        if (
            r["segment"] != b["segment"] + 1
            or s["seq"] != b["seq"]
            or not located(s, t["map"])
            or r["ip"] != "192.0.2.1"  # Redacted offline P3 samples only
            or not (
                r["tracking"]
                and not r["interrupted"]
                and r["stable"]
                and r["system_ok"]
                and r["posture"] == "站立"
                and r["imu"]
                and s["lidar"] >= 100
            )
            or s["fault"]
            or s["charging"]
            or s["version"] != "V1.6.0-17"
            or not (
                0 <= r["received"] - s["stamp"] < 1.7
                and 0 <= s["speed"] <= 0.08
                and abs(s["turn"]) <= 0.12
                and gap(s, p) <= 0.05
            )
        ):
            raise ValueError("补点缺少连续稳定的定位")
    if (
        ss[0]["stamp"] <= t["steps"][-1]["stamp"]
        or p["stamp"] != ss[-1]["stamp"]
        or any(not 0.15 <= v["stamp"] - u["stamp"] <= 1.45 for u, v in zip(ss, ss[1:]))
        or any(
            p[k] != v
            for k, v in estimate([(s["x"], s["y"], s["yaw"]) for s in ss[-6:]]).items()
        )
    ):
        raise ValueError("补点位置或时间不匹配")
    steps = t["steps"]
    ids = [q["id"] for q in steps]
    before, after = ids.index("BIKE"), ids.index("FIRE")
    i = min(range(before, after), key=lambda i: error(p, steps[i], steps[i + 1]))
    a, c = steps[i : i + 2]
    offset = error(p, a, c)
    if (
        not a["id"].startswith("V-")
        or not c["id"].startswith("V-")
        or offset > 0.85
        or abs(math.remainder(p["yaw"] - heading(a, c), 360)) > 20
        or max(gap(a, p), gap(p, c)) > 3
    ):
        raise ValueError("补点与实测轨迹或方向不匹配，须复核")
    for q in steps:
        if q["id"] in RENUMBER:
            q["original_id"] = q["id"]
            q["id"] = RENUMBER[q["id"]]
            q["label"] = {"P4": "第四处签到点，绕行后", "P5": "第五处签到点，终点前"}[
                q["id"]
            ]
    # The stored stamp is from the return trip; the chainage is an estimate only.
    ratio = (
        (p["x"] - a["x"]) * (c["x"] - a["x"]) + (p["y"] - a["y"]) * (c["y"] - a["y"])
    ) / gap(a, c) ** 2
    if not 0 < ratio < 1:
        raise ValueError("补点投影不在实测路段上")
    q = dict(
        p,
        origin="return-localized",
        distance=round(a["distance"] + ratio * (c["distance"] - a["distance"]), 3),
        distance_source="projection",
        label="第三处签到点，返程补采",
    )
    steps.insert(i + 1, q)
    if [q["id"] for q in steps if not q["id"].startswith("V-")] != ORDER5:
        raise ValueError("签到顺序不正确")
    for seg in t["segments"]:
        for key in ("from", "to"):
            seg[key] = RENUMBER.get(seg[key], seg[key])
        if seg["from"] == "BIKE":
            seg["return_stop"] = "P3"
    t.update(
        missing=["R2"],
        renumbered=RENUMBER,
        join=dict(
            point="P3",
            before=a["id"],
            after=c["id"],
            lateral_m=round(offset, 4),
            verified=False,
        ),
        note="返程补采 P3，原 P3、P4 顺延。P3 的时间戳为返程实测，里程为首程投影估计。分段统计仅反映首程。P3 进出、坡道、绕行、右转及缺测段须现场复核。",
    )
    return t


def prepare(name):
    if not name.isidentifier() or not name.startswith("Lidu_V2_"):
        raise ValueError("地图名错误")
    src = ROOT / "surveys" / f"{name}_return"
    base = ROOT / "surveys" / f"{name}_mapping"
    dest = ROOT / "surveys" / f"{name}_five"
    paths = [
        base / "points.partial",
        ROOT / "maps" / name / "mapping_poses.jsonl",
        src / "path_review.json",
        src / "P3_localized.json",
    ]
    doc, rows, original, fix = paths
    trace = review(
        json.loads(doc.read_text()),
        [json.loads(l) for l in rows.read_text().splitlines()],
    )
    if trace["map"] != name or trace != json.loads(original.read_text()):
        raise ValueError("原始轨迹校验失败")
    final = fuse(trace, json.loads(fix.read_text()))
    dest.mkdir(exist_ok=False)
    for f in paths:
        shutil.copyfile(f, dest / f.name)
    save(dest / "trial_review.json", final)
    print(dest, len(final["steps"]), final["join"])
    return dest


if __name__ == "__main__":
    import sys

    prepare(sys.argv[1])
