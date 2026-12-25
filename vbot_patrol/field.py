"""Local recorder for mapped observations. No actuation or network access."""

import json
import math
import os
import time
import tempfile
from collections import deque
from datetime import datetime
from pathlib import Path
from announcements import LINES, CHECKINS, ACCEPTED, COMPLETE, FAILED
from patrol import Patrol, number, xy, KINDS, LIMIT, export

ROOT = Path(__file__).resolve().parent


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
        f.write(
            data
            if isinstance(data, bytes)
            else json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        )
    os.replace(f.name, path)


def validate(cfg):
    Patrol(cfg)
    if not isinstance(cfg.get("name"), str) or not cfg["name"].strip():
        raise ValueError("缺少地图名")
    pts = [cfg["start"], *cfg["points"], cfg["finish"]]
    for p in pts:
        if max(map(abs, xy(p))) > 100000 or not 0 < number(p["radius"]) <= 10:
            raise ValueError("检查坐标和半径")
        if abs(number(p.get("yaw", 0))) > 180:
            raise ValueError("朝向以度为单位，范围 ±180°")
    for i, p in enumerate(pts):
        for q in pts[i + 1 :]:
            if p is pts[0] and q is pts[-1]:
                continue
            if math.dist(xy(p), xy(q)) <= p["radius"] + q["radius"]:
                raise ValueError("签到区域重叠，请核对坐标和半径")
    if (
        not 0.01 <= number(cfg["speed"]) <= 1.5
        or not 0.1 <= number(cfg["threshold"]) <= 1
    ):
        raise ValueError("需检查速度上限和识别阈值")
    return cfg


class Mission:
    def __init__(self, cfg, folder):
        self.cfg = validate(cfg)
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=False)
        save(folder / "route.json", cfg)
        self.runner = Patrol(dict(cfg, field=True))
        self.tracks = []
        self.notices = []
        self.announcements = []
        self.views = []
        self.telemetry = {}
        self.stop = ""
        self.journal = deque()
        self.evidence = {}
        self.write_after = 0
        self.last_save = -1
        self.last_frame = -1
        self.begin = time.monotonic()
        self.publish(0, True)

    def emit(self, t, op, **fields):
        row = dict(t=t, type=op, **fields)
        self.runner.feed(row)
        self.journal.append(json.dumps(row, ensure_ascii=False) + "\n")

    def snapshot(self, t, jpeg):
        if t < self.write_after:
            return
        try:
            save(self.folder / "latest.jpg", jpeg)
            self.last_frame = t
        except OSError:
            self.warn_disk(t)

    def warn_disk(self, t):
        if t >= self.write_after:
            self.runner.record(t, "warn", "存储不可用，事件缓存于内存，稍后重试")
            self.write_after = t + 2

    def flush(self):
        if self.journal:
            with (self.folder / "events.jsonl").open("a", encoding="utf-8") as f:
                f.writelines(self.journal)
            self.journal.clear()
        for name in list(self.evidence):
            save(self.folder / name, self.evidence[name])
            del self.evidence[name]

    def tick(self, t):
        if self.stop:
            return False
        if number(t) < self.runner.t:
            raise ValueError("时钟倒退")
        if t >= LIMIT:
            self.close("已到时限", LIMIT)
            return False
        self.runner.t = t
        return True

    def pose(self, t, x, y, stationary=False, arrival=None):
        """Only the navigator may supply an arrival, after stop and dwell checks."""
        if not self.tick(t):
            return
        previous_hits = len(self.runner.hits)
        self.emit(t, "pose", x=x, y=y, stationary=stationary)
        item = None
        if arrival in CHECKINS and (
            len(self.runner.hits) != previous_hits + 1
            or self.cfg["points"][previous_hits]["id"] != arrival
        ):
            raise RuntimeError("本地签到未确认，取消到点播报")
        if arrival == "END" and self.runner.finish is None:
            raise RuntimeError("签到序列不完整，取消终点播报")
        if arrival in LINES and not any(a["id"] == arrival for a in self.announcements):
            speech = LINES[arrival]
            if self.cfg.get("trial") == "lidu-5":
                if arrival in CHECKINS:
                    speech = "试跑，" + speech
                elif arrival == "END":
                    speech = "已到达终点，五个签到点已完成本地签到，本轮试跑结束。"
                elif arrival == "BIN2":
                    speech = "到达二号垃圾桶，正在检查。请及时清运垃圾，防止满溢。"
                elif arrival == "GREEN":
                    speech = "到达绿化带，正在检查。请留意黑色异物。"
            elif self.cfg.get("trial") == "lidu-4":
                if arrival == "END":
                    speech = "已到达终点，四点试跑结束。五号签到点尚未采集。"
                elif arrival in CHECKINS:
                    speech = "试跑，" + speech
            item = dict(id=arrival, speech=speech, voice="待播报", queued=t)
            self.announcements.append(item)
            self.runner.record(t, "info", arrival + " · " + item["speech"])
        # The active robot mission waits for final speech *after* braking.
        if self.runner.finish is not None and arrival != "END":
            self.close("已到终点", t)
        else:
            self.publish(t, force=item is not None)
        return item

    def observe(self, t, category, score, x, y, jpeg, frame_id, source="目标坐标"):
        cut = (
            self.cfg.get("road_threshold", self.cfg["threshold"])
            if category == KINDS[3]
            else self.cfg["threshold"]
        )
        if not self.tick(t) or number(score) < cut:
            return
        if category not in KINDS or not jpeg:
            raise ValueError("缺少异常类别或图像")
        pos = (number(x), number(y))
        # Match within each category. Multiple overlapping crops are one observation per frame.
        self.tracks = [
            a for a in self.tracks if t - a["last"] <= 2 or a.get("confirmed")
        ]
        matches = [
            a
            for a in self.tracks
            if a["category"] == category and math.dist(pos, a["xy"]) <= 3
        ]
        tr = min(matches, key=lambda a: math.dist(pos, a["xy"])) if matches else None
        if tr is None:
            self.tracks.append(
                dict(
                    category=category,
                    xy=pos,
                    first=min(t, frame_id) if type(frame_id) in (int, float) else t,
                    last=t,
                    frame=frame_id,
                    n=1,
                )
            )
            return
        if tr.get("confirmed") or frame_id == tr["frame"]:
            return
        tr.update(frame=frame_id, last=t, n=tr["n"] + 1)
        if tr["n"] < 3:
            return
        key = f"E{len(self.notices) + 1:03}"
        tr["confirmed"] = key
        self.evidence[key + ".jpg"] = jpeg
        self.emit(
            t,
            "detected",
            id=key,
            category=category,
            x=x,
            y=y,
            photo=key + ".jpg",
            first=tr["first"],
        )
        self.runner.events[key]["first"] = tr["first"]
        msg = (
            "巡检提示，"
            + dict(
                zip(
                    KINDS,
                    [
                        "垃圾桶垃圾溢出，请及时清理",
                        "自行车占用公共通道，请规范停放",
                        "绿化带内发现垃圾，请及时清理",
                        "前方道路有障碍，请注意绕行",
                        "发现模拟火情，请保持距离并通知工作人员",
                    ],
                )
            )[category]
            + "。"
        )
        if self.cfg.get("trial") == "lidu-5" and category == KINDS[4]:
            msg = "巡检演练，此处有异常火源，请保持距离并通知工作人员。"
        alarm = dict(
            id=key,
            first=tr["first"],
            kind=category,
            queued=t,
            source=source,
            speech=msg,
            voice="待播报",
            severity="高",
            score=round(score, 3),
        )
        self.notices.append(alarm)
        self.runner.record(t, "warn", key + " 高级别告警 · " + source)
        self.publish(t, True)
        return alarm

    def ack(self, t, key, ok):
        # Legacy replay/tests provide a single final acknowledgement.
        self.voice_update(key, COMPLETE if ok else FAILED, t)

    def voice_update(self, key, status, when):
        if self.stop:
            return
        item = next(a for a in self.notices + self.announcements if a["id"] == key)
        if "ended" in item:
            return
        when = max(item["queued"], number(when))
        t = max(when, self.runner.t)
        item["voice"] = status
        if status == ACCEPTED:
            item["accepted"] = when
        else:
            item["ended"] = when
        if status == COMPLETE and key in self.runner.events and t <= LIMIT:
            self.emit(t, "alert_sent", id=key)
        kind = "info" if status == ACCEPTED else "ok" if status == COMPLETE else "warn"
        self.runner.record(t, kind, key + " · " + status)
        self.publish(t, True)

    def publish(self, t, force=False):
        if not force and t - self.last_save < 0.5:
            return
        data = self.runner.report()
        data["state"] = self.stop or "记录中"
        data.update(
            notices=self.notices,
            announcements=self.announcements,
            views=self.views,
            telemetry=self.telemetry,
        )
        data["updated"] = time.time()
        data["session"] = self.folder.name
        data["frame_time"] = self.last_frame
        data["poses"] = data["poses"][-20000:]
        if t < self.write_after and not self.stop:
            return
        try:
            self.flush()
            save(self.folder / "status.json", data)
        except OSError:
            self.warn_disk(t)
        self.last_save = t

    def close(self, reason, t):
        if self.stop:
            return
        self.stop = reason
        self.runner.t = min(t, LIMIT)
        self.runner.record(self.runner.t, "info", reason)
        self.publish(self.runner.t, True)
        try:
            data = dict(
                self.runner.report(),
                state=reason,
                notices=self.notices,
                announcements=self.announcements,
                views=self.views,
                telemetry=self.telemetry,
                session=self.folder.name,
            )
            export(data, self.folder)
        except OSError:
            print("报告写入失败，请检查机载存储")


def session_name():
    return datetime.now().strftime("%Y%m%d-%H%M%S-%f")
