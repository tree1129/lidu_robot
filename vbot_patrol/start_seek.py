"""Estimate separation from the pinned V2 manual start, for display only.

No pose injection, control, mode changes or navigation decisions. The matching
limits below screen ambiguous local comparisons, not route eligibility.
"""
import contextlib
import datetime
import json
import math
import sys
import tempfile
import time
from pathlib import Path

from line_fit import DATA, NAME, cloud, move, solve
from line_review import read, sha
from receive_line import receive
from saved_track import selected
from site_survey import read_monitor
from trial_start import SITE, SITE_SHA256, PREFERENCE, PREFERENCE_SHA256
from vbot_link import IP


def validate(d, first=None):
    s = d["s"]
    if not (d["online"] and d["ip"] == IP and 0 <= d["age"] <= 1.5
            and d["tracking"] and not d["interrupted"] and d["system_ok"]
            and d["imu"] and d["posture"] == "站立" and d["stable"]):
        raise ValueError("请核对监看连接并等待大头站稳。")
    if ((s["version"], s["map"], s["keyframes"], s["seq"], s["mode"],
         s["map_status"], s["odom"]) != ("V1.6.0-17", NAME, 125, 4, 3, 4, 2)
            or s["charging"] or s["fault"] or s["lidar"] < 500
            or s["loc"] not in (0, 3)
            or not all(math.isfinite(s[k]) for k in ("stamp", "x", "y", "yaw", "speed", "turn"))
            or not 0 <= s["speed"] <= .08 or abs(s["turn"]) > .08):
        raise ValueError("请确认 V2 地图、定位状态和设备状态。")
    if first:
        if (any(d[k] != first[k] for k in ("log", "segment"))
                or s["stamp"] <= first["s"]["stamp"]):
            raise ValueError("监看会话或时间变化，本次结果已丢弃。")
        same_pose(s, first["s"])
    return s


def same_pose(s, a):
    if not (s["loc"] == a["loc"] and math.hypot(s["x"]-a["x"], s["y"]-a["y"]) <= .09
            and abs(math.remainder(s["yaw"]-a["yaw"], math.tau)) <= .06):
        raise ValueError("机位或机载定位发生变化，请停稳后重新核对。")


def reference():
    a = selected("forward")["start"]
    ref = read(PREFERENCE)
    mark = read(SITE)
    if (sha(PREFERENCE) != PREFERENCE_SHA256 or sha(SITE) != SITE_SHA256
            or ref["map"] != NAME or mark["marker"] != [a[k] for k in ("x","y","yaw")]):
        raise ValueError("起点档案已改变。")
    for side in "AB":
        file = "line_" + ref["snapshot"] + side + ".npz"
        if sha(DATA / file) != ref["hashes"][file]:
            raise ValueError("起点点云校验失败。")
    return ref, mark["marker"]


def compare(folder, tag, anchor, ref):
    poses = []
    last = anchor["stamp"]
    for side in "AB":
        for low, high, minimum in ((1.6, 4.5, .50), (.06, 1.23, .35)):
            p, rows = cloud(tag+side, low, high, 15, folder=folder)
            if low == 1.6:
                if len(rows) != 18:
                    raise ValueError("点云帧数不足。")
                for i, row in enumerate(rows):
                    s, t = row["state"], row["lidar_stamp"]
                    same_pose(s, anchor)
                    if (not 0 < t-last <= (.55 if i else 22) or row["points"] < 500
                            or not abs(t-s["stamp"]) <= .45 or s["fault"] or s["charging"]
                            or s["keyframes"] != 125 or s["version"] != anchor["version"]):
                        raise ValueError("点云时间或地图状态变化。")
                    last = t
            q, _ = cloud(ref["snapshot"]+side, low, high, 15)
            if min(len(p),len(q)) < 150:
                raise ValueError("点云覆盖不足。")
            peaks = solve(p, q, [0,0,0], radius=2.5, turn=22.5)
            best, v = peaks[0]
            if not (best >= minimum and max(abs(v[:2])) < 2.4 and abs(v[2]) < 21
                    and (len(peaks) == 1 or best - peaks[1][0] >= .08)):
                raise ValueError("与起点参考点云未得到可靠的唯一匹配。")
            poses.append([*move(v[None,:2], ref["fit"])[0], ref["fit"][2]+v[2]])
    if any(math.dist(a[:2], b[:2]) > .15 or abs(a[2]-b[2]) > 2
           for a in poses for b in poses):
        raise ValueError("两组高低层点云结果不一致，无法估算偏差。")
    return [sum(v)/len(v) for v in zip(*poses)], last


def snapshot():
    ref, marker = reference()
    first = read_monitor()
    a = validate(first)
    if a["loc"] == 3:
        pose, stamp = [a["x"], a["y"], math.degrees(a["yaw"])], a["stamp"]
        msg = "机载定位快照。请另做启动前检查。"
    else:
        anchor = dict(x=a["x"], y=a["y"], yaw=math.degrees(a["yaw"]))
        with tempfile.TemporaryDirectory(prefix="lidu-seek-") as tmp:
            for side in "AB":
                with contextlib.redirect_stdout(sys.stderr):
                    receive(Path(tmp) / ("line_" + side + ".npz"), anchor)
                validate(read_monitor(), first)
            pose, stamp = compare(Path(tmp), "", a, ref)
        msg = "与现场起点比对的估算值，不能据此导航。"
    final = validate(read_monitor(), first) if a["loc"] == 0 else a
    if not -1.5 <= final["stamp"]-stamp <= 15:
        raise ValueError("点云快照已过期。")
    return dict(ok=False, navigation=False, matched=True, loc=a["loc"], message=msg,
                distance_m=round(math.dist(pose[:2],marker[:2]),3),
                heading_error_deg=round(abs(math.remainder(pose[2]-marker[2],360)),1),
                time=datetime.datetime.fromtimestamp(stamp).strftime("%H:%M:%S"))


if __name__ == "__main__":
    try:
        result = snapshot()
    except (OSError, RuntimeError, ValueError, KeyError, SystemExit) as exc:
        message = str(exc) if isinstance(exc, ValueError) else "采样中断，请确认监看在线且机身停稳。"
        result = dict(ok=False, matched=False, navigation=False, message=message)
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
