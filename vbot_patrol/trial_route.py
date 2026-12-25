"""Measured four- or five-checkpoint field trial. Never used by the five-checkpoint contest loader."""

import hashlib
import json
import math
import re

from field import number, validate, xy
from route import angle, guard
from trial_five import ORDER5, fuse
from trial_start import MAP_NAME, REVIEW_SHA256, SEGMENT_LIMIT_M, START_RADIUS_M, preferred_position
from trial_trace import error

ORDER = "S R1 P1 P2 BIN1 BIKE FIRE ROAD PASS P3 BIN2 GREEN P4 END".split()
PIDS4 = ["P1", "P2", "P3", "P4"]


def build_trial(trace):
    five = "join" in trace
    if (
        trace.get("source") != "trial-trace-review"
        or trace.get("simulation")
        or trace.get("verified") is not False
        or not re.fullmatch(r"Lidu_V2_[A-Za-z0-9_]{1,54}", trace["map"])
        or trace["missing"] != (["R2"] if five else ["R2", "P5"])
        or type(trace["binding"]["seq"]) is not int
    ):
        raise ValueError("只接受本轮实测试跑草稿")
    raw = trace["steps"]
    ids = [p["id"] for p in raw]
    anchors = [k for k in ids if not k.startswith("V-")]
    if anchors != (ORDER5 if five else ORDER) or len(set(ids)) != len(ids):
        raise ValueError("试跑点位或顺序不匹配")
    r2 = trace["r2_candidate"]
    if not r2 or not ids.index("P4" if five else "P3") < ids.index(
        r2["id"]
    ) < ids.index("BIN2"):
        raise ValueError("缺少第二处转弯的实测轨迹")
    steps = []
    last_stamp = 0
    for i, p in enumerate(raw):
        key = p["id"]
        via = key.startswith("V-")
        if via and not re.fullmatch("V-T[0-9]{3,5}", key):
            raise ValueError("无效的轨迹点编号")
        returned = five and key == "P3"
        if (
            p["origin"]
            != ("return-localized" if returned else "trajectory" if via else "survey")
            or abs(number(p["yaw"])) > 180
            or not all(abs(v) < 100000 for v in xy(p))
        ):
            raise ValueError("点位来源或坐标不正确")
        if i and (
            not 0.35 <= math.dist(xy(raw[i - 1]), xy(p)) <= 6.001
            or last_stamp >= number(p["stamp"])
            or number(p["distance"]) < number(raw[i - 1]["distance"])
        ):
            raise ValueError("轨迹间距、时间或顺序不正确")
        if not returned:
            last_stamp = number(p["stamp"])
        steps.append(
            dict(id=key, x=p["x"], y=p["y"], yaw=p["yaw"], radius=0.22 if via else 0.28)
        )
    # Short segments must require distinct arrivals.
    for a, b in zip(steps, steps[1:]):
        r = 0.44 * math.dist(xy(a), xy(b))
        a["radius"] = min(a["radius"], r)
        b["radius"] = min(b["radius"], r)
    return validate(
        dict(
            name="丽都五点全程试跑" if five else "丽都四点全程试跑 · P5 未采集",
            trial="lidu-5" if five else "lidu-4",
            missing=[] if five else ["P5"],
            map=trace["map"],
            odom_seq=trace["binding"]["seq"],
            speed=0.38,
            command_speed=0.18,
            threshold=0.75,
            road_threshold=0.70,
            stationary_check=True,
            start=steps[0],
            finish=steps[-1],
            points=[p for p in steps if p["id"] in (PIDS4 + ["P5"] if five else PIDS4)],
            steps=steps,
            turn_candidate=r2["id"],
        )
    )


def matches(a, b):
    if type(a) is not type(b):
        return False
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(matches(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return len(a) == len(b) and all(matches(x, y) for x, y in zip(a, b))
    if isinstance(a, float):
        return math.isfinite(a) and math.isclose(a, b, abs_tol=1e-9, rel_tol=0)
    return a == b


def load_trial(path, *, historical=False):
    """Require identical build from the actual observations and the recorded path."""
    from trial_trace import review

    raw = json.loads((path / "points.partial").read_text())
    rows = [
        json.loads(l) for l in (path / "mapping_poses.jsonl").read_text().splitlines()
    ]
    trace = review(raw, rows)
    if not matches(trace, json.loads((path / "path_review.json").read_text())):
        raise ValueError("实测文件与试跑轨迹不一致")
    outbound = False
    if (path / "P3_localized.json").exists() or (path / "trial_review.json").exists():
        trace = fuse(trace, json.loads((path / "P3_localized.json").read_text()))
        proof = (path / "trial_review.json").read_bytes()
        if not matches(trace, json.loads(proof)):
            raise ValueError("补点或顺延顺序与实测文件不一致")
        outbound = hashlib.sha256(proof).hexdigest() == REVIEW_SHA256
    cfg = build_trial(trace)
    if outbound and not historical:
        if (cfg["map"], cfg["odom_seq"], cfg["trial"]) != (MAP_NAME, 4, "lidu-5"):
            raise ValueError("启动范围与实测路线不匹配")
        # S and steps[0] refer to the same point. Preserve the short-segment cap.
        a, b = cfg["steps"][:2]
        cfg["recorded_start"] = a.copy()
        # S is only a preflight reference. Navigator sends steps[1:] as before.
        a["x"], a["y"], a["yaw"] = preferred_position(a)
        if error(a, cfg["recorded_start"], b) > SEGMENT_LIMIT_M:
            raise ValueError("默认起点超出实测首段范围")
        a["radius"] = min(START_RADIUS_M, 0.44 * math.dist(xy(a), xy(b)))
        validate(cfg)
    return cfg


def validate_position(cfg, s, leg, previous=None):
    guard(s, cfg, leg is None)
    if s.get("version") != "V1.6.0-17" or s["seq"] != cfg["odom_seq"]:
        raise RuntimeError("固件或里程计参考系已改变")
    if not all(
        math.isfinite(s[k]) for k in ("stamp", "x", "y", "yaw", "speed", "turn")
    ):
        raise RuntimeError("姿态数据不完整")
    if previous and (
        not 0 <= s["stamp"] - previous["stamp"] <= 0.55
        or math.dist(xy(s), xy(previous)) > 0.35
    ):
        raise RuntimeError("位姿跳变或更新间隔过长")
    # Reject an off-route start before sending even the first goal.
    original = cfg.get("recorded_start")
    if original and leg is None and angle(s, original) > 15:
        raise RuntimeError("起点朝向与原实测路线不符")
    if leg is None and cfg["start"]["radius"] > SEGMENT_LIMIT_M:
        leg = 0
    if leg is not None:
        a, b = cfg["steps"][leg : leg + 2]
        if leg == 0 and original and error(s, original, b) > SEGMENT_LIMIT_M:
            raise RuntimeError("偏离原实测首段，停止试跑")
        if error(s, a, b) > SEGMENT_LIMIT_M:
            raise RuntimeError("偏离本段实测路线，停止试跑")
